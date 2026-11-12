#include <redox/vm.h>
/* Walk an object's resident pages in pindex order (backend iterator). */
vm_page_t vm_radix_iter_lookup_ge(struct pctrie_iter *pages, vm_pindex_t index);
vm_page_t vm_radix_iter_step(struct pctrie_iter *pages);
#define VM_RADIX_FORALL(m, pages) \
	for ((m) = vm_radix_iter_lookup_ge((pages), 0); (m) != NULL; (m) = vm_radix_iter_step(pages))
